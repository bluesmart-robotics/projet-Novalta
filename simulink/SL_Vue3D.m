classdef SL_Vue3D < matlab.System
    % Vue 3D de l'architecture : cônes de vue des capteurs du plateau et ce qu'ils voient dans
    % la scène (une trame par LiDAR, détections au niveau objet pour le radar et la caméra),
    % puis vue de côté des sites couverts. Entrée 1 : bloc « Plateau capteurs » ;
    % entrée 2 : bloc « Scène ». Calcul : sl_trace3d.

    properties (Nontunable)
        % Longueur des cônes tracés (m)
        LongueurCones = 55
        % Tracer aussi la vue de côté
        VueDeCote (1,1) logical = true
        % Enregistrer les figures en PNG (dossier simulink\figures)
        Enregistrer (1,1) logical = true
        % Nom des fichiers PNG
        NomFichier = 'architecture'
    end

    properties (Access = private)
        Fait = false
    end

    methods (Access = protected)
        function stepImpl(obj, D, S)
            if obj.Fait, return, end
            obj.Fait = true;
            A = sl_architecture(D);
            f = sl_trace3d(A, S, struct('long_cone', obj.LongueurCones, 'vue_cote', obj.VueDeCote, ...
                'enregistrer', obj.Enregistrer, 'nom', strrep(char(obj.NomFichier), '''', '')));
            for k = 1:numel(f), fprintf('Figure enregistrée : %s\n', f{k}); end
        end

        function resetImpl(obj)
            obj.Fait = false;
        end

        function n = getNumInputsImpl(~)
            n = 2;
        end

        function n = getNumOutputsImpl(~)
            n = 0;
        end

        function [n1, n2] = getInputNamesImpl(~)
            n1 = 'plateau';
            n2 = 'scène';
        end
    end

    methods (Access = protected)
        function icone = getIconImpl(~)
            icone = {'Vue 3D', 'cônes + ce que voient', 'les capteurs'};
        end
    end

    methods (Static, Access = protected)
        function header = getHeaderImpl
            header = matlab.system.display.Header('SL_Vue3D', 'Title', 'Vue 3D de l''architecture', ...
                'Text', ['Cônes de vue des capteurs du plateau et ce qu''ils voient dans la scène, ' ...
                'puis vue de côté. Lancer le modèle (Run) pour mettre à jour les figures.']);
        end

        function simMode = getSimulateUsingImpl
            simMode = 'Interpreted execution';
        end

        function flag = showSimulateUsingImpl
            flag = false;
        end
    end
end
