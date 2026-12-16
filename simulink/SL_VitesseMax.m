classdef SL_VitesseMax < matlab.System
    % Vitesse maximale sûre de l'essaim avec cette architecture : la plus grande vitesse qui
    % permet de s'arrêter avant qu'un obstacle détecté n'entre dans l'enveloppe
    % (marge + v × réaction + v² / (2 × décélération) <= portée utile). Portée utile : distance
    % à laquelle toute la section de l'enveloppe est vue à la fréquence exigée (un capteur étroit
    % ne compte que là où son champ la couvre). Entrée : bloc « Plateau capteurs ». Sortie :
    % vitesse max (km/h). Calcul : sl_bilan, figure : sl_figure_vitesse.

    properties (Nontunable)
        % Rafraîchissement exigé (Hz) — Novalta 08/12 : 5 Hz min, 10 Hz cible
        FrequenceMin = 5
        % Latence + délai avant freinage (s) — hyp. 0,2 s (Q28 : 1 s ?)
        TempsReaction = 0.2
        % Décélération de l'essaim (m/s²) — arrêt en 4 s depuis 50 km/h
        Deceleration = 3.47
        % Rayon du volume protégé autour de la charge (m) — Novalta : 10 m
        Marge = 10
        % Afficher la figure par classe d'obstacle
        AfficherFigure (1,1) logical = true
        % Enregistrer la figure en PNG (dossier simulink\figures)
        Enregistrer (1,1) logical = true
        % Nom du fichier PNG
        NomFichier = 'architecture'
    end

    properties (Access = private)
        Y = 0
        Fait = false
    end

    methods (Access = protected)
        function y = stepImpl(obj, D)
            if ~obj.Fait
                A = sl_architecture(D);
                E = exigences();
                B = sl_bilan(A, struct('f_min', obj.FrequenceMin, 't_reaction', obj.TempsReaction, ...
                    'decel', obj.Deceleration, 'marge', obj.Marge, 'dz_haut', E.H_vol/2, 'dz_bas', -E.H_vol/2));
                sl_bilan_afficher(B, 'vitesse');
                if obj.AfficherFigure
                    f = sl_figure_vitesse(B, struct('enregistrer', obj.Enregistrer, 'nom', strrep(char(obj.NomFichier), '''', '')));
                    if ~isempty(f), fprintf('Figure enregistrée : %s\n', f); end
                end
                obj.Y = 3.6 * B.vmax_globale;
                obj.Fait = true;
            end
            y = obj.Y;
        end

        function resetImpl(obj)
            obj.Fait = false;
        end

        function n = getNumInputsImpl(~)
            n = 1;
        end

        function n = getNumOutputsImpl(~)
            n = 1;
        end

        function sz = getOutputSizeImpl(~)
            sz = [1 1];
        end

        function dt = getOutputDataTypeImpl(~)
            dt = 'double';
        end

        function c = isOutputComplexImpl(~)
            c = false;
        end

        function f = isOutputFixedSizeImpl(~)
            f = true;
        end

        function n = getInputNamesImpl(~)
            n = 'plateau';
        end

        function n = getOutputNamesImpl(~)
            n = 'km/h';
        end
    end

    methods (Access = protected)
        function icone = getIconImpl(~)
            icone = {'Vitesse max sûre', 'km/h'};
        end
    end

    methods (Static, Access = protected)
        function header = getHeaderImpl
            header = matlab.system.display.Header('SL_VitesseMax', 'Title', 'Vitesse max sûre', ...
                'Text', ['Plus grande vitesse qui permet de s''arrêter avant qu''un obstacle détecté ' ...
                'n''entre dans l''enveloppe. Portée utile : section de l''enveloppe vue à la fréquence ' ...
                'exigée ; portées : catalogue (modèle objet).']);
        end

        function simMode = getSimulateUsingImpl
            simMode = 'Interpreted execution';
        end

        function flag = showSimulateUsingImpl
            flag = false;
        end
    end
end
